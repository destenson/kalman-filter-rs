# kalman_filters

[![Crates.io](https://img.shields.io/crates/v/kalman_filters.svg)](https://crates.io/crates/kalman_filters)
[![Documentation](https://docs.rs/kalman_filters/badge.svg)](https://docs.rs/kalman_filters)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

A comprehensive Kalman filter library in Rust, providing multiple filter variants for state estimation in noisy systems.

## Features

- **7 Filter Variants**: From basic linear to advanced non-linear and distributed filters
- **Generic Scalar Types**: Support for both `f32` and `f64` precision
- **Builder Pattern**: Ergonomic filter construction with dimension checks when `build()` is called
- **Numerical Stability**: The linear `KalmanFilter` uses a Joseph-form covariance update and a scale-aware Cholesky factorisation of the innovation covariance, rejects invalid or non-finite inputs, and never commits a non-finite estimate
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

## Optional Features

Enable features in your `Cargo.toml`:

```toml
[dependencies]
kalman_filters = { version = "1.0", features = ["nalgebra"] }
```

| Feature | Description |
|---------|-------------|
| `std` | Standard library support (default). The same as `std-base` plus `thread-rng` |
| `std-base` | Standard library support without `rand`'s OS random source, for targets that have none, such as `wasm32-unknown-unknown` (see [WebAssembly](#webassembly) below) |
| `thread-rng` | Unseeded particle and ensemble filters, which draw from `rand::thread_rng`. Turned on by `std` |
| `libm` | `no_std` builds: with `libm` on and `std` off, the crate builds on `core` + `alloc` and uses `libm` for float math (see [`no_std`](#no_std) below) |
| `log` | Diagnostic logging through the `log` crate (default). Without it the crate doesn't depend on `log` and every log call compiles to nothing |
| `nalgebra` | `StaticKalmanFilter` with compile-time dimensions via `nalgebra` |
| `prometheus-metrics` | Prometheus metrics for filter operations (see the `metrics_server` example) |
| `legacy` | Legacy `KalmanFilter` API compatibility layer (see the `legacy` example) |
| `adskalman` | Re-exports the `adskalman` crate for comparison |
| `tracing-subscriber` | Enhanced logging for examples |

### `no_std`

The crate can run without the standard library, on `core` + `alloc` (a global allocator is required). Turn off the default features and turn on `libm`:

```toml
[dependencies]
kalman_filters = { version = "1.1", default-features = false, features = ["libm"] }
```

Without `std`, the linear, extended, unscented, cubature, information and extended information filters, and their builders, are available. `no_std` builds need Rust 1.87 or newer, the same minimum as every other build.

These features work without `std`: `log`, `nalgebra` (including `StaticKalmanFilter`), `serde`, `adskalman`, `alloc` and `legacy`. For example:

```toml
[dependencies]
kalman_filters = { version = "1.1", default-features = false, features = ["libm", "log", "nalgebra"] }
```

These need `std`, and turn it on when enabled:

| Feature | Why it needs `std` |
|---------|--------------------|
| `parallel` | `rayon` needs operating-system threads |
| `opencv` | Binds the system OpenCV C++ libraries |
| `prometheus-metrics` | `prometheus-client` needs `std`, and the metrics use `std` timers and statics |
| `tracing-subscriber` | `tracing-subscriber` needs `std` |

The particle and ensemble filters and the distributed, consensus and sparse information filters (`HashMap` is part of their API) also need `std` or `std-base`.

Turning off the default features without turning on `libm` still builds with the standard library, with every filter available, as in 1.0.

### WebAssembly

With `std`, `rand` uses the operating system's random source through `getrandom`, which `wasm32-unknown-unknown` doesn't have, so the build fails unless the application sets up a source for `getrandom`. `std-base` gives everything `std` does without that source:

```toml
[dependencies]
kalman_filters = { version = "1.1.4", default-features = false, features = ["std-base", "log"] }
```

Without `thread-rng`, only unseeded particle and ensemble filters are missing: give their builders a `seed`, or `build()` returns `KalmanError::BuilderIncomplete("seed")`. `ParticleFilter::new` and `initialize`, and `EnsembleKalmanFilter::new` and `initialize`, which are unseeded, are not available. On targets that have an operating system, other than bare WebAssembly, unseeded filters are always available.

The following features are declared for planned work but **do not change any behavior yet** in 1.0.x:

| Feature | Planned |
|---------|---------|
| `parallel` | Parallel processing via `rayon` for ensemble/particle filters |
| `serde` | Serialization of filter state |
| `opencv` | OpenCV integration for computer vision |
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

`KalmanFilter`, `StaticKalmanFilter` and the Extended Kalman Filter use the Joseph-form covariance update, and the Unscented and Cubature filters use its sigma-point form. The Information Filter updates in information form (adding `HᵀR⁻¹H` to the information matrix), so it has no `P = (I - KH)P` step. Because `KalmanFilter::predict` returns nothing in 1.x, a predict step that would produce a non-finite estimate is skipped and logged as an error rather than reported. The Extended Kalman Filter's `predict`, the Ensemble Kalman Filter's `forecast` and the Particle Filter's `predict` do the same. The Particle Filter's `update` returns `FilterDivergence` for a NaN or infinite likelihood without changing the weights, and logs a warning when every particle has zero likelihood (the weights reset to uniform). No parallelism is implemented yet (see the `parallel` feature above).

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
