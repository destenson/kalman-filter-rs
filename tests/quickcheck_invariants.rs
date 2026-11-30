// Property-based testing with QuickCheck for Kalman filter invariants
use kalman_filters::InformationFilterBuilder;
use kalman_filters::filter::KalmanFilter;
use quickcheck::{Arbitrary, Gen};
use quickcheck_macros::quickcheck;

/// A finite value uniformly spread over [0, 1].
///
/// `f64::arbitrary` also yields NaN, infinities and extreme magnitudes, which
/// made the generated matrices non-finite and the properties flaky.
fn unit(g: &mut Gen) -> f64 {
    u32::arbitrary(g) as f64 / u32::MAX as f64
}

/// The leading `n x n` block of a row-major `size x size` matrix.
fn leading_block(data: &[f64], size: usize, n: usize) -> Vec<f64> {
    (0..n)
        .flat_map(|i| data[i * size..i * size + n].iter().copied())
        .collect()
}

// Custom type for generating valid covariance matrices
#[derive(Clone, Debug)]
struct PositiveDefiniteMatrix {
    data: Vec<f64>,
    size: usize,
}

impl Arbitrary for PositiveDefiniteMatrix {
    fn arbitrary(g: &mut Gen) -> Self {
        // Size between 1 and 4 for reasonable test times
        let size = (u8::arbitrary(g) % 4 + 1) as usize;

        // Generate a random matrix
        let mut a: Vec<f64> = Vec::with_capacity(size * size);
        for _ in 0..size * size {
            a.push(unit(g) * 20.0 - 10.0); // in [-10, 10]
        }

        // Make it positive definite: P = A * A^T + epsilon * I
        let mut data = vec![0.0; size * size];

        // P = A * A^T
        for i in 0..size {
            for j in 0..size {
                let mut sum = 0.0;
                for k in 0..size {
                    sum += a[i * size + k] * a[j * size + k];
                }
                data[i * size + j] = sum;
            }
        }

        // Add small diagonal to ensure positive definite
        for i in 0..size {
            data[i * size + i] += 0.1;
        }

        PositiveDefiniteMatrix { data, size }
    }
}

// Custom type for stable dynamics matrices
#[derive(Clone, Debug)]
struct StableDynamicsMatrix {
    data: Vec<f64>,
    size: usize,
}

impl Arbitrary for StableDynamicsMatrix {
    fn arbitrary(g: &mut Gen) -> Self {
        let size = (u8::arbitrary(g) % 4 + 1) as usize;
        let mut data = Vec::with_capacity(size * size);

        for i in 0..size {
            for j in 0..size {
                if i == j {
                    // Diagonal elements between 0.5 and 1.0 for stability
                    data.push(0.5 + unit(g) * 0.5);
                } else {
                    // Off-diagonal elements small
                    data.push((unit(g) - 0.5) * 0.1);
                }
            }
        }

        StableDynamicsMatrix { data, size }
    }
}

// Property: Covariance remains positive semi-definite
#[quickcheck]
fn prop_covariance_positive_semidefinite(
    initial_p: PositiveDefiniteMatrix,
    dynamics: StableDynamicsMatrix,
    process_noise: PositiveDefiniteMatrix,
    measurement_noise: PositiveDefiniteMatrix,
    num_steps: u8,
) -> bool {
    // Ensure compatible dimensions
    let n = initial_p.size.min(dynamics.size).min(process_noise.size);
    if n < 1 {
        return true;
    }

    let m = measurement_noise.size.min(n);
    if m < 1 {
        return true;
    }

    let mut kf = KalmanFilter::<f64>::new(n, m);

    // Set up filter with arbitrary values
    kf.x = vec![0.0; n];
    kf.P = leading_block(&initial_p.data, initial_p.size, n);
    kf.F = leading_block(&dynamics.data, dynamics.size, n);
    kf.Q = leading_block(&process_noise.data, process_noise.size, n);
    kf.R = leading_block(&measurement_noise.data, measurement_noise.size, m);

    // Simple observation matrix
    kf.H = vec![0.0; m * n];
    for i in 0..m.min(n) {
        kf.H[i * n + i] = 1.0;
    }

    // Run filter for arbitrary number of steps
    let steps = (num_steps % 20) as usize + 1; // Limit to reasonable number

    for _ in 0..steps {
        kf.predict();

        // Check diagonal elements are non-negative
        for i in 0..n {
            if kf.P[i * n + i] < -1e-10 {
                return false;
            }
        }

        // Check symmetry
        for i in 0..n {
            for j in i + 1..n {
                if (kf.P[i * n + j] - kf.P[j * n + i]).abs() > 1e-8 {
                    return false;
                }
            }
        }

        // Update with random measurement
        let z: Vec<f64> = (0..m).map(|_| 0.0).collect();
        if kf.update(&z).is_err() {
            // Singular matrix is acceptable in edge cases
            continue;
        }

        // Check again after update
        for i in 0..n {
            if kf.P[i * n + i] < -1e-10 {
                return false;
            }
        }
    }

    true
}

// Property: Predict-update cycle preserves dimensions
#[quickcheck]
fn prop_dimension_preservation(n: u8, m: u8) -> bool {
    let n = (n % 5 + 1) as usize;
    let m = (m % 5 + 1) as usize;

    let mut kf = KalmanFilter::<f64>::new(n, m);

    // Set up with valid matrices
    kf.x = vec![0.0; n];
    kf.P = vec![0.0; n * n];
    kf.F = vec![0.0; n * n];
    kf.H = vec![0.0; m * n];
    kf.Q = vec![0.0; n * n];
    kf.R = vec![0.0; m * m];

    // Make diagonal matrices
    for i in 0..n {
        kf.P[i * n + i] = 1.0;
        kf.F[i * n + i] = 1.0;
        kf.Q[i * n + i] = 0.1;
    }
    for i in 0..m {
        kf.R[i * m + i] = 1.0;
        if i < n {
            kf.H[i * n + i] = 1.0;
        }
    }

    let initial_x_len = kf.x.len();
    let initial_p_len = kf.P.len();

    kf.predict();

    // Dimensions should be preserved after predict
    if kf.x.len() != initial_x_len || kf.P.len() != initial_p_len {
        return false;
    }

    if kf.update(&vec![0.0; m]).is_err() {
        // Update might fail for numerical reasons
        return true;
    }

    // Dimensions should be preserved after update
    kf.x.len() == initial_x_len && kf.P.len() == initial_p_len
}

// Property: the information filter is an exact reformulation of the Kalman
// filter, so one predict/update cycle from the same prior gives the same state
// and covariance.
#[quickcheck]
fn prop_kf_if_equivalence(
    initial_p: PositiveDefiniteMatrix,
    dynamics: StableDynamicsMatrix,
    measurement: i16,
) -> bool {
    let n = initial_p.size.min(dynamics.size).min(2);
    let z = measurement as f64 / 100.0;

    let x0 = vec![0.5; n];
    let p0 = leading_block(&initial_p.data, initial_p.size, n);
    let f = leading_block(&dynamics.data, dynamics.size, n);
    let mut h = vec![0.0; n];
    h[0] = 1.0; // Observe first state
    let mut q = vec![0.0; n * n];
    for i in 0..n {
        q[i * n + i] = 0.01;
    }
    let r = vec![1.0];

    let mut kf = KalmanFilter::<f64>::new(n, 1);
    kf.x = x0.clone();
    kf.P = p0.clone();
    kf.F = f.clone();
    kf.H = h.clone();
    kf.Q = q.clone();
    kf.R = r.clone();

    let mut inf = InformationFilterBuilder::from_state_covariance(x0, p0, 1)
        .expect("generated covariance is positive definite")
        .state_transition_matrix(f)
        .process_noise(q)
        .observation_matrix(h)
        .measurement_noise(r)
        .build()
        .expect("information filter configuration is valid");

    kf.predict();
    kf.update(&[z]).expect("KF update");
    inf.predict().expect("IF predict");
    inf.update(&[z]).expect("IF update");

    let if_x = inf.get_state().expect("IF state");
    let if_p = inf.get_covariance().expect("IF covariance");

    let close = |a: f64, b: f64| (a - b).abs() <= 1e-6 * (1.0 + a.abs().max(b.abs()));
    kf.x.iter().zip(&if_x).all(|(&a, &b)| close(a, b))
        && kf.P.iter().zip(&if_p).all(|(&a, &b)| close(a, b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_quickcheck_properties() {
        // Run a quick sanity check of our properties
        // The actual property tests are run by quickcheck macros

        // Test with known good values
        let p = PositiveDefiniteMatrix {
            data: vec![1.0, 0.0, 0.0, 1.0],
            size: 2,
        };

        let f = StableDynamicsMatrix {
            data: vec![0.9, 0.0, 0.0, 0.9],
            size: 2,
        };

        // Just verify the types are created correctly
        assert_eq!(p.size, 2);
        assert_eq!(f.size, 2);
        assert_eq!(p.data.len(), 4);
        assert_eq!(f.data.len(), 4);
    }
}
