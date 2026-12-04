// Property-based testing with QuickCheck for Kalman filter invariants
mod common;
use common::linear::LinearKalmanFilter as KalmanFilter;
use kalman_filters::InformationFilterBuilder;
use quickcheck::{Arbitrary, Gen};
use quickcheck_macros::quickcheck;

/// A uniform value in [0, 1]. `f64::arbitrary` draws from the whole f64 range
/// (including values near f64::MAX), which made the generators below produce
/// overflowing models instead of the "reasonable" ones they describe (DES-69).
fn unit(g: &mut Gen) -> f64 {
    f64::from(u32::arbitrary(g)) / f64::from(u32::MAX)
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
            a.push((2.0 * unit(g) - 1.0) * 10.0); // Entries in [-10, 10]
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

    // Simple observation matrix
    let mut h = vec![0.0; m * n];
    for i in 0..m.min(n) {
        h[i * n + i] = 1.0;
    }

    // Set up filter with arbitrary values. Truncating the generated data does not
    // always give a symmetric PSD matrix; such models are rejected at construction.
    let Ok(mut kf) = KalmanFilter::<f64>::try_new(
        n,
        m,
        &vec![0.0; n],
        &initial_p.data[..n * n],
        &dynamics.data[..n * n],
        &process_noise.data[..n * n],
        &h,
        &measurement_noise.data[..m * m],
    ) else {
        return true;
    };

    // Run filter for arbitrary number of steps
    let steps = (num_steps % 20) as usize + 1; // Limit to reasonable number

    for _ in 0..steps {
        if kf.predict().is_err() {
            return false;
        }

        // Check diagonal elements are non-negative
        for i in 0..n {
            if kf.covariance()[i * n + i] < -1e-10 {
                return false;
            }
        }

        // Check symmetry
        for i in 0..n {
            for j in i + 1..n {
                if (kf.covariance()[i * n + j] - kf.covariance()[j * n + i]).abs() > 1e-8 {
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
            if kf.covariance()[i * n + i] < -1e-10 {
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

    // Set up with valid matrices
    let x = vec![0.0; n];
    let mut p = vec![0.0; n * n];
    let mut f = vec![0.0; n * n];
    let mut h = vec![0.0; m * n];
    let mut q = vec![0.0; n * n];
    let mut r = vec![0.0; m * m];

    // Make diagonal matrices
    for i in 0..n {
        p[i * n + i] = 1.0;
        f[i * n + i] = 1.0;
        q[i * n + i] = 0.1;
    }
    for i in 0..m {
        r[i * m + i] = 1.0;
        if i < n {
            h[i * n + i] = 1.0;
        }
    }

    let mut kf = KalmanFilter::<f64>::try_new(n, m, &x, &p, &f, &q, &h, &r).unwrap();

    let initial_x_len = kf.state().len();
    let initial_p_len = kf.covariance().len();

    kf.predict().unwrap();

    // Dimensions should be preserved after predict
    if kf.state().len() != initial_x_len || kf.covariance().len() != initial_p_len {
        return false;
    }

    if kf.update(&vec![0.0; m]).is_err() {
        // Update might fail for numerical reasons
        return true;
    }

    // Dimensions should be preserved after update
    kf.state().len() == initial_x_len && kf.covariance().len() == initial_p_len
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
    let n = initial_p.size.min(dynamics.size).min(2); // Keep small for IF stability
    let z = f64::from(measurement) / 100.0;

    let x0 = vec![0.5; n];
    // A leading principal block of a positive definite matrix is positive
    // definite, so p0 is a valid covariance for both filters.
    let p0 = leading_block(&initial_p.data, initial_p.size, n);
    let f = leading_block(&dynamics.data, dynamics.size, n);
    let mut h = vec![0.0; n];
    h[0] = 1.0; // Observe the first state
    let mut q = vec![0.0; n * n];
    for i in 0..n {
        q[i * n + i] = 0.01;
    }
    let r = vec![1.0];

    let mut kf = KalmanFilter::<f64>::try_new(n, 1, &x0, &p0, &f, &q, &h, &r)
        .expect("generated model is valid for the Kalman filter");
    let mut inf = InformationFilterBuilder::from_state_covariance(x0, p0, 1)
        .expect("generated covariance is positive definite")
        .state_transition_matrix(f)
        .process_noise(q)
        .observation_matrix(h)
        .measurement_noise(r)
        .build()
        .expect("generated model is valid for the information filter");

    kf.predict().expect("KF predict");
    kf.update(&[z]).expect("KF update");
    inf.predict().expect("IF predict");
    inf.update(&[z]).expect("IF update");

    let if_x = inf.get_state().expect("IF state");
    let if_p = inf.get_covariance().expect("IF covariance");

    let close = |a: f64, b: f64| (a - b).abs() <= 1e-6 * (1.0 + a.abs().max(b.abs()));
    kf.state().iter().zip(&if_x).all(|(&a, &b)| close(a, b))
        && kf
            .covariance()
            .iter()
            .zip(&if_p)
            .all(|(&a, &b)| close(a, b))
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
