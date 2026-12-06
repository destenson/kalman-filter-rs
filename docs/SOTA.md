# State of the Art Review: Kalman Filter Implementations

## Executive Summary

This document compares `kalman_filters` with other Kalman filter implementations: first with the other Rust crates, then with the leading libraries in Python, C, C++, Java, Julia, MATLAB and R. Where a library could be run, it was benchmarked with the same model and sizes on one of two machines. Each set of tables names its machine and includes `kalman_filters` measured on that machine, so ratios are only compared within one machine. Everything else is marked as not measured.

Last updated 2026-12-06, for `kalman_filters` 1.1.1.

### Key Findings

- `kalman_filters` has the widest range of filter types of any general-purpose crate: KF, EKF, UKF, CKF, information (including extended, sparse and distributed/consensus forms), ensemble and particle filters. No other crate in the survey covers CKF, EnKF and distributed information filtering together.
- It is behind the state of the art in four areas:
  - **Speed.** On the linear and extended filters it is 3 to 9 times slower than the fastest crate, and about 1.7 to 1.9 times slower than smelly's dynamically sized filters, which have the same kind of runtime-sized API. Its UKF is closer: 1.7 times slower than the fastest at n = 32, and faster there than kfilter, typed-kalman and smelly's static UKF.
  - **Static sizes.** Only the linear filter has a statically sized form (`StaticKalmanFilter`, behind the `nalgebra` feature), and it is no faster than the `Vec`-based filter. Most competitors are built on const generics or nalgebra's generic dimensions throughout.
  - **Smoothers and numerically robust forms.** It has no RTS or fixed-lag smoother, and no square-root or UD form. adskalman, kalmanfilt, minikalman, typed-kalman and bayes_estimate each have at least one of these.
  - **Embedded.** The crate builds for `no_std` targets but needs a global allocator, and the particle and ensemble filters need `std`. minikalman, typed-kalman, kfilter and adskalman run without an allocator.
- The `serde` feature exists, but in 1.1.1 no type implements `Serialize` or `Deserialize`. Among the main crates below, only kfilter has working serde support.
- Against other languages, the fastest C and C++ libraries (mherb/kalman, TinyEKF) are in the same range as the fastest Rust crates, and 1.2 to 11 times faster than `kalman_filters`. OpenCV's linear filter is slower than ours at n = 4 and 12 but faster at n = 32; Apache Commons Math's is slower at every size. FilterPy in Python is 27 to 64 times slower than ours at n = 4, but its linear filter and EKF are faster than ours at n = 32, where NumPy's matrix products dominate.
- In features, FilterPy, LowLevelParticleFilters.jl and MATLAB's tracking filters offer what `kalman_filters` lacks: smoothers, IMM, and (FilterPy and LowLevelParticleFilters.jl) square-root forms, alongside ensemble or particle filters.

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


## Other Languages

### Libraries compared

The libraries below were chosen as the most used or most complete general-purpose Kalman filter libraries in each language. Versions and dates are from each project's package registry or repository on 2026-12-06.

| Library | Language | Version (date) | KF | EKF | UKF | CKF | Information | Square-root | EnKF | Particle | Smoother | Other | License |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **kalman_filters** | Rust | 1.1.1 (2026-12) | ✅ | ✅ | ✅ | ✅ | ✅ | ❌ | ✅ | ✅ | ❌ | distributed and sparse information filters | MIT |
| [FilterPy] | Python | 2.0.0 (2026-10) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | ◐ resampling helpers only | ✅ RTS, fixed-lag | IMM, MMAE, fading memory, H∞, g-h, least squares, discrete Bayes | MIT |
| [pykalman] | Python | 0.11.2 (2026-01) | ✅ | ❌ | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ | EM parameter learning | BSD |
| [dynamax] | Python (JAX) | 1.0.3 (2026-10) | ✅ | ✅ | ✅ | not checked | not checked | not checked | ❌ | ❌ | ✅ | HMMs, EM, SGD and HMC parameter estimation | MIT |
| [OpenCV] `cv::KalmanFilter` | C++ | 4.x (4.6.0 measured) | ✅ | ◐ the user updates the matrices | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | | Apache-2.0 |
| [mherb/kalman] | C++ (Eigen, header-only) | no releases; last commit 2018-08 | ◐ via the EKF | ✅ | ✅ | ❌ | ❌ | ✅ square-root EKF and UKF | ❌ | ❌ | ❌ | compile-time sizes | MIT |
| [TinyEKF] | C (single header) | no releases; last commit 2026-04 | ◐ via the EKF | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | no heap, compile-time sizes, float or double, for microcontrollers | MIT |
| [Apache Commons Math] | Java | 3.6.1 (2016) | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | | Apache-2.0 |
| [LowLevelParticleFilters.jl] | Julia | not checked | ✅ | ✅ (automatic Jacobians) | ✅ | not listed | not listed | ✅ square-root KF and EKF | ✅ | ✅ several kinds | ✅ Kalman and particle smoothers | iterated EKF, IMM, Rao-Blackwellized PF (experimental) | not checked |
| MATLAB [Sensor Fusion and Tracking Toolbox] | MATLAB | proprietary | ✅ | ✅ | ✅ | ✅ | not listed | not listed | not listed | ✅ | ✅ fixed-interval and fixed-lag (since R2021a) | alpha-beta, IMM, Gaussian-sum, PHD filters | proprietary |
| [KFAS] | R | 1.6.0 (2025-05) | ✅ | not listed | not listed | not listed | not listed | not listed | not listed | not listed | ✅ | non-Gaussian (exponential-family) observations | GPL-2 or later |

✅ yes, ◐ partly, ❌ no, "not listed": not in the project's documentation as read for this review. FilterPy, pykalman and the C, C++ and Java libraries were checked against their installed or downloaded source. The other rows come from each project's documentation and were not run here.

### Performance

#### Setup

- Same model, sizes and machine as the Rust benchmarks above: constant velocity, n = 4, 12 and 32, Q = 10⁻³·I, R = 0.1·I, P₀ = I, dt = 0.1, every measurement 1.0, f64 throughout, and UKF parameters α = 0.1, β = 2, κ = 0. One iteration is one predict and one update.
- Timing outside Rust: a 0.5 s warm-up (2 s for Java), then 40 samples of about 50 ms each; the cell is the median time per iteration, and the mean of two runs. For Java it is the median of four JVM runs, because the first run was up to 1.9 times slower. The Rust cells are the criterion means from the tables above. The two methods agree closely for steady loops like these, but they are not identical.
- Toolchains: g++ 13.3 with `-O3 -DNDEBUG` and no `-march=native` (Rust was also built for generic x86-64), Eigen 3.4.0, OpenCV 4.6.0 (Ubuntu package), mherb/kalman at commit 9f40c2f, TinyEKF at commit ba0d2a9, Python 3.13 with NumPy 2.5.3 (OpenBLAS 0.3.34), FilterPy 2.0.0, pykalman 0.11.2, OpenJDK 21.0.13 with commons-math3 3.6.1.
- The EKF rows of mherb/kalman and TinyEKF also serve as their linear filters, because neither has a separate linear KF.
- Agreement check: after 200 steps of the same measurement sequence, OpenCV, mherb/kalman (EKF and UKF), TinyEKF, FilterPy (KF, EKF and UKF), pykalman and Commons Math all end with the same state as the Rust crates, to six significant digits, and the same covariance, except mherb/kalman's UKF. Its covariance is larger by exactly Q, which suggests it adds the process noise at a different point in the cycle.

#### Results

Time per predict + update, lower is better. The factor in brackets is relative to the fastest library in that column, across all languages.

#### Linear Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 553 ns (8.9×) | 3.72 µs (3.1×) | 41.9 µs (3.2×) |
| Fastest Rust crate | 62 ns, kfilter (fastest) | 1.19 µs, smelly static (fastest) | 13.0 µs, smelly dynamic (fastest) |
| OpenCV `cv::KalmanFilter` (C++) | 2.56 µs (40.9×) | 4.54 µs (3.8×) | 28.6 µs (2.2×) |
| Apache Commons Math (Java) | 1.79 µs (28.7×) | 10.3 µs (8.7×) | 96.2 µs (7.4×) |
| FilterPy (Python) | 15.2 µs (244×) | 17.0 µs (14.2×) | 30.6 µs (2.4×) |
| pykalman (Python) | 219 µs (3501×) | 220 µs (185×) | 233 µs (18.0×) |

#### Extended Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 595 ns (9.0×) | 3.73 µs (3.0×) | 42.3 µs (3.2×) |
| Fastest Rust crate | 71 ns, kfilter (1.1×) | 1.23 µs, smelly static (fastest) | 13.0 µs, smelly dynamic (fastest) |
| mherb/kalman (C++, Eigen) | 66 ns (fastest) | 2.81 µs (2.3×) | 35.4 µs (2.7×) |
| TinyEKF (C) | 86 ns (1.3×) | 1.25 µs (1.0×) | 36.4 µs (2.8×) |
| FilterPy (Python) | 18.0 µs (273×) | 19.1 µs (15.6×) | 29.4 µs (2.3×) |

#### Unscented Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 1.68 µs (10.7×) | 8.75 µs (2.6×) | 73.9 µs (1.7×) |
| Fastest Rust crate | 308 ns, smelly static (2.0×) | 3.91 µs, kfilter (1.2×) | 43.3 µs, smelly dynamic (fastest) |
| mherb/kalman (C++, Eigen) | 157 ns (fastest) | 3.36 µs (fastest) | 43.9 µs (1.0×) |
| FilterPy (Python) | 107 µs (680×) | 214 µs (63.7×) | 528 µs (12.2×) |

#### Julia, Octave and R, measured on a workstation

These were measured on a different machine from every table above, so they get their own tables. The reference row is `kalman_filters` re-run on the same machine with the same timing loop, and the factor in brackets is relative to it: below 1× means faster than `kalman_filters`.

- Machine: AMD Ryzen Threadripper PRO 3955WX (16 cores), x86-64 Linux. Every process was pinned to one core with `taskset`, and the BLAS libraries of Julia and Octave were limited to one thread.
- Model, sizes, f64 and UKF parameters as in the setup above. Timing: a 0.5 s warm-up, then 40 samples of about 50 ms each; the cell is the median time per iteration, and the mean of two runs. The two runs agreed within 5% on every cell.
- Reference: `kalman_filters` 1.1.1 from crates.io with default features, Rust 1.97.1, timed by a plain loop with the same warm-up and sampling instead of criterion.
- Julia 1.13.4 with [LowLevelParticleFilters.jl] 3.40.0 and StaticArrays 1.9.26, calling `predict!` then `correct!`. It was run twice: with ordinary `Matrix` arrays, and with `SMatrix` static arrays (sizes fixed at compile time) at n = 4 and 12. Static arrays were not run at n = 32, where StaticArrays' own guidance is to use ordinary arrays. The EKF is given constant Jacobian functions, so no automatic differentiation is timed. Its linear update is `(I − KH)P`, symmetrised, and each update also computes the measurement log-likelihood.
- LowLevelParticleFilters.jl 3.40.0's UKF throws at n = 12 and 32 with these parameters: for more than 8 states, with a negative centre weight (which α = 0.1 gives), its covariance routine scales an immutable static matrix in place. The UKF cells at n = 12 and 32 pass a copy of the library's own covariance routine with only that product made mutable, through the filter's `state_cov` and `cov` options.
- GNU Octave 8.4.0. Octave's control package only designs steady-state gains (`kalman`, `dlqe`), so the Octave rows are a hand-written predict and update loop, not a library: Cholesky-based gain, `(I − KH)P` symmetrised for the KF and EKF, and `P − KSKᵀ` for the UKF. They show what a straightforward Octave script costs, not what MATLAB's tracking filters cost.
- R 4.3.3 with [FKF] 0.2.6, [KFAS] 1.6.0 and [dlm] 1.1.6.1, linear filter only; none of them offers an EKF or UKF. All three filter a whole series per call and have no single predict-and-update step, so each sample times one call over 200 measurements and the cell is that time divided by 200. KFAS was called through `KFS` with smoothing off.
- Agreement check: after 200 steps, every Julia, Octave and R filter ends with the same state and covariance as `kalman_filters` to six significant digits.

Linear Kalman filter:

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 1.02 µs | 4.76 µs | 59.9 µs |
| LowLevelParticleFilters.jl, static arrays (Julia) | 206 ns (0.20×) | 1.54 µs (0.32×) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 2.41 µs (2.4×) | 5.17 µs (1.1×) | 25.9 µs (0.43×) |
| FKF (R, per step of a 200-step call) | 1.78 µs (1.8×) | 4.01 µs (0.84×) | 19.3 µs (0.32×) |
| KFAS (R, per step of a 200-step call) | 3.30 µs (3.2×) | 6.58 µs (1.4×) | 30.1 µs (0.50×) |
| dlm (R, per step of a 200-step call) | 7.42 µs (7.3×) | 37.2 µs (7.8×) | 274 µs (4.6×) |
| Hand-written loop (Octave) | 39.6 µs (39×) | 47.3 µs (9.9×) | 69.7 µs (1.2×) |

Extended Kalman filter:

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 1.08 µs | 5.23 µs | 63.0 µs |
| LowLevelParticleFilters.jl, static arrays (Julia) | 264 ns (0.24×) | 2.40 µs (0.46×) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 2.36 µs (2.2×) | 5.27 µs (1.0×) | 27.4 µs (0.43×) |
| Hand-written loop (Octave) | 47.7 µs (44×) | 56.5 µs (11×) | 79.6 µs (1.3×) |

Unscented Kalman filter:

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 2.49 µs | 11.1 µs | 90.3 µs |
| LowLevelParticleFilters.jl, static arrays (Julia) | 554 ns (0.22×) | 11.1 µs (1.0×) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 1.48 µs (0.59×) | 13.9 µs (1.2×) | 70.7 µs (0.78×) |
| Hand-written loop (Octave) | 91.5 µs (37×) | 116 µs (10×) | 166 µs (1.8×) |

On this machine `kalman_filters` itself took between 1.2 and 1.8 times as long as on the virtual machine above, so absolute times from the two sets of tables should not be compared.

#### Not measured

- MATLAB: needs a licence, so it was not run.
- dynamax: not run. It targets JAX's compiled, batched inference, so timing single predict and update steps from Python would not reflect how it is meant to be used.
- R: no EKF or UKF was timed, because none of the R packages above offers one.
- FilterPy's CKF, EnKF, information and square-root filters, and every smoother: not timed.

#### Reading the numbers

- mherb/kalman and TinyEKF use compile-time sizes and the `P − KHP` covariance update, like the fastest Rust crates, and land in the same range.
- OpenCV and Commons Math allocate matrices in every call, so their fixed overhead dominates at small sizes. Python libraries pay roughly 15 µs of interpreter and NumPy overhead per step, which is why FilterPy is slow at n = 4 but competitive at n = 32.
- Only pykalman's step-by-step `filter_update` was timed; its batch `filter` method over a whole sequence was not.

## Our Rust Implementation Innovations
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
5. ✅ Publish benchmarks vs competitors in Rust, C, C++, Java, Python, Julia, Octave and R (MATLAB not run: needs a licence)

### Success Metrics
- Become the most downloaded Kalman filter crate on crates.io
- Achieve 1000+ GitHub stars within 12 months
- Get adopted by 3+ major robotics/autonomous projects
- Maintain <5% performance overhead vs C++
- Zero safety issues reported

---
*Document Version: 1.2.0*  
*Last Updated: 2026-12-06*  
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

[FilterPy]: https://pypi.org/project/filterpy/
[pykalman]: https://pypi.org/project/pykalman/
[dynamax]: https://github.com/probml/dynamax
[OpenCV]: https://docs.opencv.org/4.x/dd/d6a/classcv_1_1KalmanFilter.html
[mherb/kalman]: https://github.com/mherb/kalman
[TinyEKF]: https://github.com/simondlevy/TinyEKF
[Apache Commons Math]: https://commons.apache.org/proper/commons-math/
[LowLevelParticleFilters.jl]: https://github.com/baggepinnen/LowLevelParticleFilters.jl
[Sensor Fusion and Tracking Toolbox]: https://www.mathworks.com/help/fusion/
[KFAS]: https://cran.r-project.org/package=KFAS
[FKF]: https://cran.r-project.org/package=FKF
[dlm]: https://cran.r-project.org/package=dlm
