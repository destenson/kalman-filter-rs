# kalman_filters

[![Crates.io](https://img.shields.io/crates/v/kalman_filters.svg)](https://crates.io/crates/kalman_filters)
[![Documentation](https://docs.rs/kalman_filters/badge.svg)](https://docs.rs/kalman_filters)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

A comprehensive Kalman filter library in Rust, providing multiple filter variants for state estimation in noisy systems.

## Features

- **7 Filter Variants**: From basic linear to advanced non-linear and distributed filters
- **Generic Scalar Types**: Support for both `f32` and `f64` precision
- **Builder Pattern**: Ergonomic filter construction with dimension checks when `build()` is called
- **Numerical Stability**: The linear `KalmanFilter` uses a Joseph-form covariance update (with the default `stable-update` feature) and a scale-aware Cholesky factorisation of the innovation covariance, rejects invalid or non-finite inputs at construction, and with the `strict` feature rejects non-finite measurements and never commits a non-finite estimate
- **Logging Support**: Built-in diagnostics via the `log` crate
- **Optional Features**: Static matrices via `nalgebra`, Prometheus metrics, and more

## Filter Variants

### Linear Filters
- **Kalman Filter (KF)**: Standard linear filter for systems with Gaussian noise
- **Information Filter (IF)**: Dual form using information matrix (inverse covariance)

### Non-linear Filters
- **Extended Kalman Filter (EKF)**: Linearization via Jacobians for non-linear systems
- **Unscented Kalman Filter (UKF)**: Sigma point sampling for better non-linear handling
- **Cubature Kalman Filter (CKF)**: High-dimensional non-linear estimation

### Advanced Filters
- **Ensemble Kalman Filter (EnKF)**: Monte Carlo approach with ensemble members
- **Particle Filter (PF)**: Sequential Monte Carlo for non-Gaussian distributions

## Quick Start

Add to your `Cargo.toml`:

```toml
[dependencies]
kalman_filters = "1"
```

### Basic Example

```rust
use kalman_filters::KalmanFilterBuilder;

// Create a 2D position/velocity tracker
let mut kf = KalmanFilterBuilder::new(2, 1)  // 2 states, 1 measurement
    .initial_state(vec![0.0, 0.0])            // position, velocity
    .initial_covariance(vec![
        1.0, 0.0,
        0.0, 1.0,
    ])
    .transition_matrix(vec![
        1.0, 0.1,  // position += velocity * dt
        0.0, 1.0,  // velocity unchanged
    ])
    .process_noise(vec![
        0.001, 0.0,
        0.0,   0.001,
    ])
    .observation_matrix(vec![1.0, 0.0])       // measure position only
    .measurement_noise(vec![0.1])
    .build()
    .unwrap();

// Prediction step
kf.predict();

// Update with measurement
kf.update(&[1.5]).unwrap();

let state = kf.state();
println!("Position: {:.2}, Velocity: {:.2}", state[0], state[1]);
```

### Non-linear Example (EKF)

```rust
use kalman_filters::{ExtendedKalmanFilter, NonlinearSystem};

// Define your non-linear system
struct PendulumSystem {
    g: f64,  // gravity
    l: f64,  // length
}

impl NonlinearSystem<f64> for PendulumSystem {
    fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
        let theta = state[0];
        let theta_dot = state[1];
        vec![
            theta + theta_dot * dt,
            theta_dot - (self.g / self.l) * theta.sin() * dt,
        ]
    }
    
    fn measurement(&self, state: &[f64]) -> Vec<f64> {
        vec![state[0]]  // measure angle only
    }
    
    fn state_jacobian(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
        let theta = state[0];
        vec![
            1.0, dt,
            -(self.g / self.l) * theta.cos() * dt, 1.0,
        ]
    }
    
    fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
        vec![1.0, 0.0]
    }
    
    fn state_dim(&self) -> usize { 2 }
    fn measurement_dim(&self) -> usize { 1 }
}

// Use the EKF
let system = PendulumSystem { g: 9.81, l: 1.0 };
let mut ekf = ExtendedKalmanFilter::new(
    system,
    vec![0.1, 0.0],        // initial state
    vec![0.01, 0.0, 0.0, 0.01],  // initial covariance
    vec![0.001, 0.0, 0.0, 0.001], // process noise
    vec![0.01],            // measurement noise
    0.01,                  // dt
).unwrap();

ekf.predict();
ekf.update(&[0.09]).unwrap();
```

## Time step per call

The nonlinear filters store the time step `dt` they pass to the model. For irregular sampling, `predict_dt(dt)` runs one predict with a different step and leaves the stored `dt` unchanged. It is on `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `CubatureKalmanFilter` and `ExtendedInformationFilter`, as `predict_dt(motion_model, dt)` on `ParticleFilter`, and as `forecast_dt(dt)` on `EnsembleKalmanFilter`; with the `parallel` feature each one that has a `_par` step also has `predict_dt_par` or `forecast_dt_par`. The process noise is used as stored, so when it depends on the time step, set it before the call. A `dt` that is not finite and greater than zero returns `KalmanError::InvalidParameter` and leaves the filter unchanged.

The linear `KalmanFilter`, `StaticKalmanFilter` and `InformationFilter` have no `predict_dt`: their time step is built into the transition matrix `F` and the process noise `Q`, so change those instead.

## Update safeguards

`KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter` choose the safeguards of `update` with `UpdateOptions`. Which preset is the default depends on the `stable-update` feature, which is in the default features:

| Build | Default update |
|-------|----------------|
| Default features, or any build with `stable-update` | `UpdateOptions::checked()`: Joseph-form covariance update, and an update whose covariance is not PSD to working precision is refused |
| `default-features = false` without `stable-update` | `UpdateOptions::fast()`: `P = P - K(HP)` and no PSD check. Cheaper, but on ill-conditioned models the covariance can become indefinite without an error |

To keep the checked default when you turn off the default features, add the feature:

```toml
kalman_filters = { version = "1.2", default-features = false, features = ["std", "stable-update"] }
```

To choose a preset whatever the features, set it on the builder (`update_options(UpdateOptions::fast())`), on `StaticKalmanFilter` with `with_update_options(..)`, or for one call with `update_with(measurement, options)`. Cargo features are additive, so if any crate in your dependency graph turns `stable-update` on, every user of this crate in that build gets the checked default. With the `strict` feature a non-finite measurement or result is rejected whichever preset is used.

## Optional Features

Enable features in your `Cargo.toml`:

```toml
[dependencies]
kalman_filters = { version = "1.0", features = ["nalgebra"] }
```

| Feature | Description |
|---------|-------------|
| `std` | Standard library support (default) |
| `rand` | The particle and ensemble filters, their builders and `FilterRng`: everything in the crate that draws random numbers (default). Without it the crate doesn't depend on `rand` or `rand_distr` |
| `stable-update` | The default update is `UpdateOptions::checked()`, the Joseph-form covariance update with a PSD check (default). Without it the default is `UpdateOptions::fast()`; see [Update safeguards](#update-safeguards) |
| `strict` | Per-step finiteness checks: `update` rejects a non-finite measurement, and predict and update refuse to commit a non-finite state or covariance (the step returns an error, or for a predict that cannot return one, is skipped and logged). Off by default; without it those values are committed |
| `small-dims` | Copies of the predict and update kernels specialised to each small size: state dimension n up to 7 for `f64` and 9 for `f32`, any measurement dimension m up to n. Predict + update of `KalmanFilter` and `ExtendedKalmanFilter` is 30-55% faster at those sizes, with identical results, for about 270 KB more code for `f64` and 320 KB (Cortex-M) to 500 KB (x86_64) for `f32`, per scalar type used. Other sizes are unaffected |
| `libm` | `no_std` builds: with `libm` on and `std` off, the crate builds on `core` + `alloc` and uses `libm` for float math (see [`no_std`](#no_std) below) |
| `log` | Diagnostic logging through the `log` crate (default). Without it the crate doesn't depend on `log` and every log call compiles to nothing |
| `nalgebra` | `StaticKalmanFilter` with compile-time dimensions via `nalgebra` |
| `prometheus-metrics` | Prometheus metrics for filter operations (see the `metrics_server` example) |
| `chacha` | `seed_chacha(u64)` on the particle and ensemble filter builders: a seed that gives the same results across `rand` releases (see `seed(u64)`). Turns on `rand` |
| `adskalman` | Re-exports the `adskalman` crate for comparison |
| `tracing-subscriber` | Enhanced logging for examples |
| `parallel` | `_par` versions of the particle, ensemble, unscented and cubature filter steps that run on `rayon`'s thread pool (see [Parallel processing](#parallel-processing)) |

### `no_std`

The crate can run without the standard library, on `core` + `alloc` (a global allocator is required). Turn off the default features and turn on `libm`, and `stable-update` to keep the checked default update (see [Update safeguards](#update-safeguards)):

```toml
[dependencies]
kalman_filters = { version = "1.2", default-features = false, features = ["libm", "stable-update"] }
```

Leave out `stable-update` to make `UpdateOptions::fast()` the default update.

Without `std`, the linear, extended, unscented, cubature, information and extended information filters, and their builders, are available. `no_std` builds need Rust 1.87 or newer, the same minimum as every other build.

These features work without `std`: `stable-update`, `strict`, `small-dims`, `log`, `nalgebra` (including `StaticKalmanFilter`), `serde`, `adskalman` and `alloc`. For example:

```toml
[dependencies]
kalman_filters = { version = "1.2", default-features = false, features = ["libm", "stable-update", "log", "nalgebra"] }
```

#### Microcontrollers

CI builds the `no_std` configuration, with `libm` alone, with each `no_std` feature on its own and with all of them together, on stable and on Rust 1.87, for these targets:

| Target | Example boards |
|--------|----------------|
| `thumbv7em-none-eabihf` | Cortex-M4F / M7: Arduino Nano 33 BLE, Arduino Portenta H7, STM32F4 |
| `thumbv6m-none-eabi` | Cortex-M0+: Arduino Zero, Arduino Nano RP2040 Connect, Raspberry Pi Pico |
| `riscv32imc-unknown-none-elf` | ESP32-C3 |
| `riscv32imac-unknown-none-elf` | ESP32-C6, ESP32-H2 |
| `wasm32-unknown-unknown` | Bare WebAssembly |

CI also runs the same builds for the Xtensa chips, with Espressif's Xtensa Rust toolchain (installed by [`espup`](https://github.com/esp-rs/espup)) and `-Zbuild-std=core,alloc`:

| Target | Example boards |
|--------|----------------|
| `xtensa-esp32-none-elf` | ESP32 |
| `xtensa-esp32s2-none-elf` | ESP32-S2 |
| `xtensa-esp32s3-none-elf` | ESP32-S3 |

```sh
espup install --targets esp32,esp32s2,esp32s3
cargo +esp build -Zbuild-std=core,alloc --no-default-features --features libm,stable-update --target xtensa-esp32-none-elf
```

CI only builds for these targets; nothing is run on hardware. Your firmware has to provide the global allocator, for example `embedded-alloc` on Cortex-M or `esp-alloc` on ESP32. 8-bit AVR boards such as the Arduino Uno, Nano and Mega are not supported: they have 2 to 8 KB of RAM, and the filters allocate on the heap.

These need `std`, and turn it on when enabled:

| Feature | Why it needs `std` |
|---------|--------------------|
| `parallel` | `rayon` needs operating-system threads |
| `chacha` | It only applies to the particle and ensemble filters, which need `std` |
| `opencv` | Binds the system OpenCV C++ libraries |
| `prometheus-metrics` | `prometheus-client` needs `std`, and the metrics use `std` timers and statics |
| `tracing-subscriber` | `tracing-subscriber` needs `std` |

The `opencv` feature works with any `opencv` crate from 0.88.4 to 0.102, and uses the one your application already depends on. opencv 0.99 and newer need Rust 1.88; with Rust 1.87, depend on `opencv` 0.98 or older.

The particle and ensemble filters (they need the `rand` feature and draw from `rand`'s thread RNG, which needs operating-system entropy) and the distributed, consensus and sparse information filters (`HashMap` is part of their API) also need `std`.

Turning off the default features without turning on `libm` still builds with the standard library, with every filter available as in 1.0 except the particle and ensemble filters, which need the `rand` feature.

The following features are declared for planned work but **do not change any behavior yet** in 1.0.x:

| Feature | Planned |
|---------|---------|
| `serde` | Serialization of filter state |
| `alloc` | Allocation-only (no `std`) builds |

## Advanced Usage

### Information Filter for Sensor Networks

```rust
use kalman_filters::information::DistributedInformationFilter;

// Distributed information filter over a 2-state system
let mut network = DistributedInformationFilter::<f64>::new(2);

// Add sensor nodes with an initial information matrix Y and vector y
network.add_node(0, vec![1.0, 0.0, 0.0, 1.0], vec![0.0, 0.0]).unwrap();
network.add_node(1, vec![1.0, 0.0, 0.0, 1.0], vec![0.0, 0.0]).unwrap();

// Connect nodes 0 and 1 with a communication delay of 1 step
network.connect_nodes(0, 1, 1).unwrap();

// Node 0 observes the first state component
network
    .local_update(0, &[1.0], &[1.0, 0.0], &[0.1])
    .unwrap();

// Exchange information between nodes
network.process_messages().unwrap();

let consensus = network.get_consensus_state().unwrap();
println!("Consensus state: {:?}", consensus);
```

See `examples/if_sensor_network.rs` for a full sensor network simulation.

### Particle Filter for Non-Gaussian Systems

```rust
use kalman_filters::{ParticleFilterBuilder, ResamplingStrategy};

let mut pf = ParticleFilterBuilder::<f64>::new(2, 1000) // 2 states, 1000 particles
    .initial_mean(vec![0.0, 1.0])
    .initial_std(vec![0.5, 0.5])
    .process_noise_std(vec![0.1, 0.1])
    .measurement_noise_std(vec![0.1])
    .dt(0.1)
    .resampling_strategy(ResamplingStrategy::Systematic)
    .build()
    .unwrap();

// Predict with custom dynamics: f(state, dt) -> new state
pf.predict(|state, dt| vec![state[0] + state[1] * dt, state[1]]);

// Update with a measurement and a likelihood function: f(state, measurement) -> likelihood
pf.update(&[0.1], |state, measurement| {
    let err = measurement[0] - state[0];
    (-0.5 * err * err / 0.01).exp()
})
.unwrap();

let estimate = pf.mean();
println!("Estimate: {:?}", estimate);
```

## Logging and Diagnostics

The library uses the `log` crate for diagnostics. Enable logging with any `log` backend, for example `env_logger` (add it to your own dependencies):

```rust,ignore
use log::info;
env_logger::init();

// Your filter operations will now log diagnostic information
info!("Starting Kalman filter estimation");
```

Set log level via environment variable:
```bash
RUST_LOG=debug cargo run
```

## Performance

The library is optimized for:
- **Cache efficiency**: Row-major matrix storage
- **Numerical stability**: Joseph-form update and exact covariance symmetry in the linear and extended filters, condition checking
- **Zero-cost abstractions**: Generic programming with monomorphization

`KalmanFilter`, `StaticKalmanFilter` and the Extended Kalman Filter use the Joseph-form covariance update by default (see [Update safeguards](#update-safeguards)), and the Unscented and Cubature filters use its sigma-point form. The Information Filter updates in information form (adding `HᵀR⁻¹H` to the information matrix), so it has no `P = (I - KH)P` step. Because `KalmanFilter::predict` returns nothing in 1.x, a predict step that would produce a non-finite estimate is skipped and logged as an error rather than reported. In 2.x, `KalmanFilter::predict` returns a `Result`, so callers can detect and handle this case. The Extended Kalman Filter's `predict`, the Ensemble Kalman Filter's `forecast` and the Particle Filter's `predict` do the same. The Particle Filter's `update` returns `FilterDivergence` for a NaN or infinite likelihood without changing the weights, and logs a warning when every particle has zero likelihood (the weights reset to uniform). The `_par` methods of the `parallel` feature handle these cases in the same way.

### Parallel processing

With the `parallel` feature, these methods can run the per-particle, per-member or per-point work on `rayon`'s thread pool. The serial methods are unchanged:

| Filter | Parallel methods | What runs in parallel |
|--------|------------------|-----------------------|
| `ParticleFilter` | `predict_par`, `update_par`, `update_gaussian_par` | The motion model and process noise, and the likelihoods |
| `EnsembleKalmanFilter` | `forecast_par`, `update_par`, `update_localized_par` | The state transition and measurement function of each member, the ensemble covariances and the member updates |
| `UnscentedKalmanFilter`, `CubatureKalmanFilter` | `predict_par`, `update_par` | The state transition and measurement function of each sigma or cubature point |

The closures and systems they call must be `Sync`. Each method gives the same result as its serial counterpart, except that `ParticleFilter::predict_par` draws its process noise from each thread's own random number generator, so its draws differ (with the same distribution).

Threads only pay off when a step has enough work to cover the cost of handing it to the pool, so each `_par` method decides for itself whether to use them. Every filter with `_par` methods has a `parallel_tuning` field (a `ParallelTuning`) that times each of its `_par` steps:

- The first call of a step runs serially. If it took longer than the budget, the next call runs on the pool, and from then on the step uses whichever of its last serial and parallel runs was faster. Every 64th call measures both again, so the choice follows changes in your model's cost.
- The default budget is `2 * overhead * p / (p - 1)`, where `p` is the number of threads in rayon's pool and `overhead` is the cost of one hand-off to it, measured once per process in well under a millisecond. With one thread the `_par` methods always run serially.
- To set the budget yourself, use `parallel_budget(..)` on the builder or `ParallelTuning::set_budget`.

So calling the `_par` methods is never much slower than calling the serial ones, and is faster when the work is large. Measured on a 4-core cloud VM, where the default budget came to about 175 µs (serial time / `_par` time, above 1 is faster):

| Workload | Speedup |
|----------|---------|
| Particle filter predict, 4 states, O(n) motion model: 1,000 / 10,000 / 100,000 particles | 0.98 / 0.98 / 1.27 |
| Particle filter predict, motion model of about 0.5 µs per call: 100 / 1,000 / 10,000 / 100,000 particles | 1.00 / 1.77 / 2.18 / 3.02 |
| Particle filter Gaussian update: 1,000 / 10,000 / 100,000 particles | 1.01 / 0.99 / 1.57 |
| Ensemble forecast, n = 12, model of about 1.6 µs per call: 50 / 100 / 500 / 2,000 members | 0.99 / 1.01 / 2.02 / 2.69 |
| Ensemble update, n = 32: 100 / 500 / 2,000 members | 0.98 / 1.28 / 1.75 |
| Unscented or cubature predict + update, n = 4 / 12 / 32, O(n) model | 0.87 / 0.97 / 1.00 |

Without the switching, the same `_par` calls ran as slowly as 0.02 to 0.6 times serial speed for the small workloads in this table. The remaining cost at the smallest sizes is the timing itself, a fraction of a microsecond per call.

## Examples

Run the examples:

```bash
# Simple 1D tracking
cargo run --example simple_1d

# Sensor network with Information Filter
cargo run --example if_sensor_network

# Logging demonstration
RUST_LOG=debug cargo run --example logging_demo
```

## Documentation

Full API documentation is available at [docs.rs/kalman_filters](https://docs.rs/kalman_filters).

## Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## Acknowledgments

This library was originally created in a weekend with Claude Code. Special thanks to all contributors and the Rust scientific computing community.
