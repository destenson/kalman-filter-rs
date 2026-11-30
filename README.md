# kalman_filters

[![Crates.io](https://img.shields.io/crates/v/kalman_filters.svg)](https://crates.io/crates/kalman_filters)
[![Documentation](https://docs.rs/kalman_filters/badge.svg)](https://docs.rs/kalman_filters)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

A comprehensive Kalman filter library in Rust, providing multiple filter variants for state estimation in noisy systems.

## Features

- **7 Filter Variants**: From basic linear to advanced non-linear and distributed filters
- **Generic Scalar Types**: Support for both `f32` and `f64` precision
- **Builders**: one builder per filter variant; configuration is validated when `build()` runs
- **Covariance symmetrization**: the linear and extended filters re-symmetrize the covariance after each update
- **Logging Support**: Built-in diagnostics via the `log` crate
- **Optional Features**: fixed-size filters via `nalgebra` and Prometheus metrics; see [Optional Features](#optional-features)

## Filter Variants

### Linear Filters
- **Kalman Filter (KF)**: Standard linear filter for systems with Gaussian noise
- **Information Filter (IF)**: Dual form using information matrix (inverse covariance)

### Non-linear Filters
- **Extended Kalman Filter (EKF)**: Linearization via Jacobians for non-linear systems
- **Unscented Kalman Filter (UKF)**: Sigma point sampling for better non-linear handling
- **Cubature Kalman Filter (CKF)**: Spherical-radial cubature rule instead of tuned sigma points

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
use kalman_filters::{KalmanFilterBuilder, KalmanFilterTrait};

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
use kalman_filters::{ExtendedKalmanFilterBuilder, NonlinearSystem};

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
let mut ekf = ExtendedKalmanFilterBuilder::new(system)
    .initial_state(vec![0.1, 0.0])
    .initial_covariance(vec![0.01, 0.0, 0.0, 0.01])
    .process_noise(vec![0.001, 0.0, 0.0, 0.001])
    .measurement_noise(vec![0.01])
    .dt(0.01)
    .build()
    .unwrap();

ekf.predict();
ekf.update(&[0.09]).unwrap();
```

## Optional Features

Enable features in your `Cargo.toml`:

```toml
[dependencies]
kalman_filters = { version = "1", features = ["nalgebra"] }
```

| Feature | Description |
|---------|-------------|
| `std` | Standard library support (default) |
| `naive-matrix` | Pure Rust matrix backend (default, and currently the only selectable `matrix::DefaultBackend`) |
| `nalgebra` | Adds `StaticKalmanFilter`, a filter with compile-time dimensions. `KalmanFilterBuilder::build()` then returns it, backed by nalgebra matrices, for (states, measurements) of (1,1), (2,1), (3,1), (4,2) and (6,3). It does not change `matrix::DefaultBackend`; see [docs/BLAS_SETUP.md](docs/BLAS_SETUP.md) |
| `prometheus-metrics` | Prometheus counters and timers for filter operations (`kalman_filters::metrics`) |
| `tracing-subscriber` | Pulls in `tracing-subscriber` for the examples' log output |
| `serde`, `parallel`, `opencv` | Only enable the optional dependency. No code in the crate uses them yet |
| `blas-backend`, `openblas-system`, `openblas-static` | ndarray/OpenBLAS backend, which does not build yet; see [docs/BLAS_SETUP.md](docs/BLAS_SETUP.md) |

## Advanced Usage

### Information Filter for Sensor Networks

```rust
use kalman_filters::information::DistributedInformationFilter;

// Two nodes estimating a 2-state system, starting from weak prior information
let mut network = DistributedInformationFilter::<f64>::new(2);
let prior_y = vec![0.1, 0.0, 0.0, 0.1]; // information matrix Y = P^-1
let prior_v = vec![0.0, 0.0];           // information vector y = Y x
network.add_node(0, prior_y.clone(), prior_v.clone()).unwrap();
network.add_node(1, prior_y, prior_v).unwrap();
network.connect_nodes(0, 1, 0).unwrap(); // no communication delay

// Each node measures one state; the update is shared with its neighbours
network.local_update(0, &[1.0], &[1.0, 0.0], &[0.1]).unwrap();
network.local_update(1, &[2.0], &[0.0, 1.0], &[0.1]).unwrap();
network.process_messages().unwrap();

let consensus = network.get_consensus_state().unwrap();
println!("Consensus state: {:?}", consensus);
```

### Particle Filter for Non-Gaussian Systems

```rust
use kalman_filters::{ParticleFilterBuilder, ResamplingStrategy};

let mut pf = ParticleFilterBuilder::<f64>::new(2, 1000) // 2 states, 1000 particles
    .initial_mean(vec![0.0, 0.0])
    .initial_std(vec![1.0, 1.0])
    .process_noise_std(vec![0.1, 0.1])
    .measurement_noise_std(vec![0.1])
    .dt(0.1)
    .resampling_strategy(ResamplingStrategy::Systematic)
    .build()
    .unwrap();

// Predict with custom dynamics: (state, dt) -> next state
pf.predict(|state, dt| vec![state[0] + state[1] * dt, state[1] * 0.9]);

// Update with a likelihood function: (state, measurement) -> likelihood
pf.update(&[1.0], |state, z| {
    let residual = z[0] - state[0];
    (-0.5 * residual * residual / 0.01).exp()
})
.unwrap();

println!("Estimated mean: {:?}", pf.mean());
```

## Logging and Diagnostics

The library uses the `log` crate for diagnostics. Enable logging to see filter operations:

```rust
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

The dynamically sized filters store matrices as row-major `Vec<T>`; with the `nalgebra` feature, the builder returns a nalgebra-backed `StaticKalmanFilter` for the dimensions listed above. The covariance update uses the simple form `P = (I - K H) P` followed by symmetrization, not the Joseph form. No benchmark comparing backends or other libraries has been recorded yet, so this README makes no speed claims. `cargo bench` runs the benchmarks in `benches/kalman_benchmarks.rs`.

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
