# State of the Art Review: Kalman Filter Implementations

## Executive Summary

This document compares `kalman_filters` with other Kalman filter implementations: first with the other Rust crates, then with widely used libraries in Python, C, C++, Java, Julia, MATLAB and R. Where a library could be run, it was benchmarked with the same model and sizes on the same machine; everything else is marked as not measured.

Last updated 2026-12-06, for `kalman_filters` 1.1.1.

### Key Findings

- `kalman_filters` has the widest range of filter types of any general-purpose crate: KF, EKF, UKF, CKF, information (including extended, sparse and distributed/consensus forms), ensemble and particle filters. No other crate in the survey covers CKF, EnKF and distributed information filtering together.
- It is behind the state of the art in four areas:
  - **Speed.** On the linear and extended filters it is 2.7 to 13 times slower than the fastest crate, and 1.5 to 3.2 times slower than smelly's dynamically sized filters, which have the same kind of runtime-sized API. Its UKF is closer: 1.6 times slower than the fastest at n = 32, and faster there than kfilter, typed-kalman and smelly's static UKF.
  - **Static sizes.** Only the linear filter has a statically sized form (`StaticKalmanFilter`, behind the `nalgebra` feature), and it is faster than the `Vec`-based filter only at small sizes: 1.8 times at n = 4, and no faster at n = 32. Most competitors are built on const generics or nalgebra's generic dimensions throughout.
  - **Smoothers and numerically robust forms.** It has no RTS or fixed-lag smoother, and no square-root or UD form. adskalman, kalmanfilt, minikalman, typed-kalman and bayes_estimate each have at least one of these.
  - **Embedded.** The crate builds for `no_std` targets but needs a global allocator, and the particle and ensemble filters need `std`. minikalman, typed-kalman, kfilter and adskalman run without an allocator.
- The `serde` feature exists, but in 1.1.1 no type implements `Serialize` or `Deserialize`. Among the main crates below, only kfilter has working serde support.
- Against other languages, the fastest C and C++ libraries (mherb/kalman, TinyEKF) are in the same range as the fastest Rust crates, and 1.1 to 14 times faster than `kalman_filters`. OpenCV's linear filter is slower than ours at n = 4 and 12 but faster at n = 32; Apache Commons Math's is slower at every size. FilterPy in Python is 30 to 78 times slower than ours at n = 4, but its linear filter and EKF are faster than ours at n = 32, where NumPy's matrix products dominate. LowLevelParticleFilters.jl with static arrays is 3.7 to 4.4 times faster than ours at n = 4, and FKF in R is 2.9 times faster on the linear filter at n = 32.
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

- One iteration is one predict step and one update step, measured with criterion 0.7 (500 ms warm-up, 2 s measurement, 40 samples). Each table cell is the mean of two full runs; the two runs agreed within 5% on all but five cells, the largest difference being 16% (minikalman at n = 4).
- Model: constant velocity with `axes` independent axes, state `[p0, v0, p1, v1, …]` with n = 2·axes, positions measured (m = n/2). Q = 10⁻³·I, R = 0.1·I, P₀ = I, dt = 0.1, every measurement component 1.0. Sizes: n = 4, 12 and 32.
- EKF: the same linear model passed as a nonlinear model with constant Jacobians, so it measures each crate's EKF overhead. UKF: Merwe scaled sigma points with α = 0.1, β = 2, κ = 0, and the process and measurement functions passed as closures or model types.
- f64 throughout. Bench profile, Rust 1.97.1, x86-64 Linux, on an AMD Ryzen Threadripper PRO 3955WX (16 cores), with every benchmark process pinned to one core with `taskset`. Absolute times will differ on other machines; the ratios are what matter.
- Versions: kalman_filters 1.1.1 (with the `nalgebra` feature for `StaticKalmanFilter`), smelly 0.2.0, adskalman 0.18.0, kfilter 0.5.1, typed-kalman 0.1.1, minikalman 0.9.1 (`std` feature; filters built with its `alloc` builders, so the fixed-size buffers sit on the heap).
- Agreement check: after 200 steps of the same measurement sequence, the linear filters of kalman_filters (both forms), smelly, kfilter, typed-kalman and minikalman, and the UKFs of kalman_filters and smelly, all end with the same state and covariance to six significant digits. adskalman and the other EKF and UKF implementations were not part of that check.

#### Results

Time per predict + update, lower is better. The factor in brackets is relative to the fastest crate in that column.

##### Linear Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 904 ns (13×) | 4.65 µs (2.8×) | 56.0 µs (3.2×) |
| **kalman_filters** `StaticKalmanFilter` | 509 ns (7.3×) | 4.26 µs (2.5×) | 58.1 µs (3.3×) |
| smelly (dynamic) | 541 ns (7.8×) | 3.14 µs (1.9×) | 17.8 µs (fastest) |
| smelly (static) | 116 ns (1.7×) | 1.67 µs (fastest) | 25.0 µs (1.4×) |
| adskalman | 140 ns (2.0×) | 2.93 µs (1.7×) | 42.2 µs (2.4×) |
| kfilter | 69 ns (fastest) | 2.08 µs (1.2×) | 31.3 µs (1.8×) |
| typed-kalman | 140 ns (2.0×) | 3.20 µs (1.9×) | 44.4 µs (2.5×) |
| minikalman | 170 ns (2.4×) | 2.75 µs (1.6×) | 38.0 µs (2.1×) |

##### Extended Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 986 ns (11×) | 4.65 µs (2.7×) | 56.1 µs (3.2×) |
| smelly (dynamic) | 560 ns (6.3×) | 3.05 µs (1.8×) | 17.7 µs (fastest) |
| smelly (static) | 120 ns (1.3×) | 1.71 µs (fastest) | 25.4 µs (1.4×) |
| kfilter | 89 ns (fastest) | 2.28 µs (1.3×) | 33.1 µs (1.9×) |
| typed-kalman | 142 ns (1.6×) | 3.22 µs (1.9×) | 43.9 µs (2.5×) |

##### Unscented Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 2.45 µs (6.9×) | 11.0 µs (2.0×) | 90.5 µs (1.6×) |
| smelly (dynamic) | 1.50 µs (4.2×) | 7.07 µs (1.3×) | 55.4 µs (fastest) |
| smelly (static) | 408 ns (1.1×) | 5.97 µs (1.1×) | 118 µs (2.1×) |
| kfilter | 357 ns (fastest) | 5.61 µs (fastest) | 116 µs (2.1×) |
| typed-kalman | 367 ns (1.0×) | 8.57 µs (1.5×) | 169 µs (3.0×) |

#### Not measured

- adskalman and minikalman EKF and UKF, bayes_estimate, kalmanfilt and every crate in "Other crates found": not benchmarked. adskalman has no UKF and leaves EKF linearization to the caller; minikalman's EKF and UKF and bayes_estimate need model code that was not written for this comparison.
- Information, cubature, ensemble and particle filters: no comparable implementation of the same model was benchmarked, so there are no numbers for them.
- f32, embedded targets, code size and memory use: not measured. minikalman publishes Cortex-M instruction counts and typed-kalman states a Cortex-M4F image under 14 KB; neither claim was checked here.

#### Reading the numbers

- The crates do not all do the same arithmetic. kalman_filters, adskalman, typed-kalman and minikalman use the Joseph-form covariance update by default. smelly and kfilter use the shorter `P − KHP` form and then symmetrize P, which costs fewer matrix products. kfilter also inverts the innovation covariance explicitly, where the others factor it.
- At n = 32 the dynamically sized filters (smelly dynamic, and kalman_filters for the UKF) beat the statically sized ones. The cause was not profiled for this comparison; large static matrices are copied on the stack, and nalgebra uses different matrix-product code for dynamic sizes.
- kalman_filters' `Vec` API does its own linear algebra and allocates new vectors and matrices in every predict and update step, which dominates at small sizes. Its `StaticKalmanFilter` takes about half the time at n = 4 but stays more than 4 times slower than smelly's static filter.

### Where kalman_filters stands

Ahead:

- Breadth of filter types: CKF, ensemble filtering with localization, and sparse and distributed information filtering are not offered together by any other general-purpose crate in the survey.
- Built-in logging and, behind the `prometheus-metrics` feature, Prometheus metrics; no other crate in the survey exports metrics.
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

- Same model, sizes and machine as the Rust benchmarks above: constant velocity, n = 4, 12 and 32, Q = 10⁻³·I, R = 0.1·I, P₀ = I, dt = 0.1, every measurement 1.0, f64 throughout, and UKF parameters α = 0.1, β = 2, κ = 0. One iteration is one predict and one update. Every process was pinned to one core, and the BLAS libraries of Python, Julia and Octave were limited to one thread.
- Timing outside Rust: a 0.5 s warm-up (2 s for Java), then 40 samples of about 50 ms each; the cell is the median time per iteration, and the mean of two runs, which agreed within 5% on every cell. For Java it is the median of four JVM runs, because single JVM runs vary more. The Rust cells are the criterion means from the tables above. The two methods agree closely for steady loops like these, but they are not identical: timing `kalman_filters` with the same loop as the other languages gives times between equal and 13% higher than criterion.
- Toolchains: g++ 13.3 with `-O3 -DNDEBUG` and no `-march=native` (Rust was also built for generic x86-64), Eigen 3.4.0, OpenCV 4.6.0 (Ubuntu package), mherb/kalman at commit 9f40c2f, TinyEKF at commit ba0d2a9, Python 3.13.9 with NumPy 2.5.3 (OpenBLAS 0.3.34), FilterPy 2.0.0, pykalman 0.11.2, OpenJDK 21.0.13 with commons-math3 3.6.1, Julia 1.13.4 with [LowLevelParticleFilters.jl] 3.40.0 and StaticArrays 1.9.26, GNU Octave 8.4.0, and R 4.3.3 with [FKF] 0.2.6, [KFAS] 1.6.0 and [dlm] 1.1.6.1.
- The EKF rows of mherb/kalman and TinyEKF also serve as their linear filters, because neither has a separate linear KF.
- LowLevelParticleFilters.jl is called with `predict!` then `correct!`. It was run with ordinary `Matrix` arrays and with `SMatrix` static arrays (sizes fixed at compile time); static arrays were not run at n = 32, where StaticArrays' own guidance is to use ordinary arrays. The EKF is given constant Jacobian functions, so no automatic differentiation is timed. Its linear update is `(I − KH)P`, symmetrised, and each update also computes the measurement log-likelihood.
- LowLevelParticleFilters.jl 3.40.0's UKF throws at n = 12 and 32 with these parameters: for more than 8 states, with a negative centre weight (which α = 0.1 gives), its covariance routine scales an immutable static matrix in place. The UKF cells at n = 12 and 32 pass a copy of the library's own covariance routine with only that product made mutable, through the filter's `state_cov` and `cov` options.
- Octave's control package only designs steady-state gains (`kalman`, `dlqe`), so the Octave rows are a hand-written predict and update loop, not a library: Cholesky-based gain, `(I − KH)P` symmetrised for the KF and EKF, and `P − KSKᵀ` for the UKF. They show what a straightforward Octave script costs, not what MATLAB's tracking filters cost.
- FKF, KFAS and dlm offer only the linear filter, and all three filter a whole series per call with no single predict-and-update step. Each sample times one call over 200 measurements, and the cell is that time divided by 200. KFAS was called through `KFS` with smoothing off.
- Agreement check: after 200 steps of the same measurement sequence, OpenCV, mherb/kalman (EKF and UKF), TinyEKF, FilterPy (KF, EKF and UKF), pykalman, Commons Math, LowLevelParticleFilters.jl (every row), the Octave loops, FKF, KFAS and dlm all end with the same state as the Rust crates, to six significant digits, and the same covariance, except mherb/kalman's UKF. Its covariance is larger by exactly Q, which suggests it adds the process noise at a different point in the cycle.

#### Results

Time per predict + update, lower is better. The factor in brackets is relative to the fastest library in that column, across all languages.

#### Linear Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 904 ns (13×) | 4.65 µs (3.0×) | 56.0 µs (3.2×) |
| Fastest Rust crate | 69 ns, kfilter (fastest) | 1.67 µs, smelly static (1.1×) | 17.8 µs, smelly dynamic (fastest) |
| OpenCV `cv::KalmanFilter` (C++) | 3.65 µs (53×) | 5.87 µs (3.8×) | 35.1 µs (2.0×) |
| Apache Commons Math (Java) | 3.03 µs (44×) | 20.8 µs (14×) | 287 µs (16×) |
| FilterPy (Python) | 27.6 µs (398×) | 32.2 µs (21×) | 52.0 µs (2.9×) |
| pykalman (Python) | 329 µs (4747×) | 334 µs (217×) | 350 µs (20×) |
| LowLevelParticleFilters.jl, static arrays (Julia) | 206 ns (3.0×) | 1.54 µs (fastest) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 2.41 µs (35×) | 5.17 µs (3.4×) | 25.9 µs (1.5×) |
| FKF (R, per step of a 200-step call) | 1.78 µs (26×) | 4.01 µs (2.6×) | 19.3 µs (1.1×) |
| KFAS (R, per step of a 200-step call) | 3.30 µs (48×) | 6.58 µs (4.3×) | 30.1 µs (1.7×) |
| dlm (R, per step of a 200-step call) | 7.42 µs (107×) | 37.2 µs (24×) | 274 µs (15×) |
| Hand-written loop (Octave) | 39.6 µs (572×) | 47.3 µs (31×) | 69.7 µs (3.9×) |

#### Extended Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 986 ns (14×) | 4.65 µs (2.7×) | 56.1 µs (3.2×) |
| Fastest Rust crate | 89 ns, kfilter (1.3×) | 1.71 µs, smelly static (fastest) | 17.7 µs, smelly dynamic (fastest) |
| mherb/kalman (C++, Eigen) | 71 ns (fastest) | 3.77 µs (2.2×) | 39.0 µs (2.2×) |
| TinyEKF (C) | 89 ns (1.3×) | 1.79 µs (1.0×) | 49.2 µs (2.8×) |
| FilterPy (Python) | 33.8 µs (477×) | 37.7 µs (22×) | 53.6 µs (3.0×) |
| LowLevelParticleFilters.jl, static arrays (Julia) | 264 ns (3.7×) | 2.40 µs (1.4×) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 2.36 µs (33×) | 5.27 µs (3.1×) | 27.4 µs (1.6×) |
| Hand-written loop (Octave) | 47.7 µs (673×) | 56.5 µs (33×) | 79.6 µs (4.5×) |

#### Unscented Kalman filter

| Library | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** 1.1.1 (Rust) | 2.45 µs (12×) | 11.0 µs (2.4×) | 90.5 µs (1.9×) |
| Fastest Rust crate | 357 ns, kfilter (1.7×) | 5.61 µs, kfilter (1.2×) | 55.4 µs, smelly dynamic (1.1×) |
| mherb/kalman (C++, Eigen) | 211 ns (fastest) | 4.55 µs (fastest) | 48.2 µs (fastest) |
| FilterPy (Python) | 191 µs (908×) | 393 µs (86×) | 970 µs (20×) |
| LowLevelParticleFilters.jl, static arrays (Julia) | 554 ns (2.6×) | 11.1 µs (2.4×) | not run |
| LowLevelParticleFilters.jl, ordinary arrays (Julia) | 1.48 µs (7.0×) | 13.9 µs (3.0×) | 70.7 µs (1.5×) |
| Hand-written loop (Octave) | 91.5 µs (434×) | 116 µs (25×) | 166 µs (3.4×) |

#### Not measured

- MATLAB: needs a licence, so it was not run.
- dynamax: not run. It targets JAX's compiled, batched inference, so timing single predict and update steps from Python would not reflect how it is meant to be used.
- R: no EKF or UKF was timed, because none of the R packages above offers one.
- FilterPy's CKF, EnKF, information and square-root filters, and every smoother: not timed.

#### Reading the numbers

- mherb/kalman and TinyEKF use compile-time sizes and the `P − KHP` covariance update, like the fastest Rust crates, and land in the same range.
- OpenCV and Commons Math allocate matrices in every call, so their fixed overhead dominates at small sizes. Python libraries pay roughly 25 to 35 µs of interpreter and NumPy overhead per step on this machine, which is why FilterPy is slow at n = 4 but competitive at n = 32.
- Only pykalman's step-by-step `filter_update` was timed; its batch `filter` method over a whole sequence was not.

## Practices in other libraries

Practices seen in the Kalman filter libraries of other languages that apply to a Rust crate.

### MATLAB
- An example for each filter type.
- Sensor-fusion examples that combine IMU, GPS and vision measurements.
- Tools that tune the noise parameters automatically.

### C++
- Matrix sizes fixed at compile time through templates, so the size checks cost nothing at run time.
- Vectorized (SIMD) matrix operations.
- Predictable memory use: no allocation during predict and update.

### Python
- Documentation that teaches the theory alongside the API.
- Plotting and debugging tools for inspecting a filter run.
- Standard test datasets for examples and tests.

### Julia
- One API shared by every filter type, through multiple dispatch.
- Jacobians computed by automatic differentiation.
- Filters that can be used from probabilistic-programming tools.

## Conclusion

`kalman_filters` has the widest range of filter types among the Rust crates surveyed. It is behind the best Rust crates in speed, statically sized and allocation-free filters, smoothers, and square-root forms; the measured comparison above shows by how much.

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
